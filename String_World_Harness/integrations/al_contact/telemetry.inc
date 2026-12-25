// Included inside ContactSystem::Impl. Native arrays are downloaded, never written.
// The Python adapter evaluates -gradient(E_incremental)/dt^2. lambda is kept RAW.
    bool observation_enabled = false;
    std::vector<unsigned char> observation_fr_types;
    int observation_pairs = 0;
    double observation_mu = 0;
    DeviceArray<unsigned char> observation_type;
    DeviceArray<int4> observation_idx;
    DeviceArray<real3> observation_grad, observation_x;
    DeviceArray<real> observation_q, observation_lambda, observation_gap, observation_coeff;

    void capture_observation(const real3* xh, const real3* xa) {
        observation_pairs=n_pairs;
        observation_mu=double(params.mu);
        const int limit=std::getenv("H4D_AL_MAX_CONTACTS") ? std::atoi(std::getenv("H4D_AL_MAX_CONTACTS")) : 4096;
        if(n_pairs+n_fr>limit) return;
        observation_type.copy_from(type); observation_idx.copy_from(idx);
        observation_grad.copy_from(grad4); observation_lambda.copy_from(lambda);
        observation_gap.copy_from(gap); observation_coeff.copy_from(coeff);
        observation_q.resize(std::max(1,n_pairs)); observation_x.resize(sb.n_vertices);
        CS_CUDA_CHECK(cudaMemcpy(observation_x.data(),xh,size_t(sb.n_vertices)*sizeof(real3),cudaMemcpyDeviceToDevice));
        if(n_pairs) {
            k_pair_scalar_grad<<<grid_for(n_pairs),kBlock>>>(n_pairs,idx.data(),gap_folded.data(),grad4.data(),
                coeff.data(),xh,xa,observation_q.data());
            CS_CUDA_KERNEL_CHECK();
        }
    }

    void observe_friction_types() {
        observation_fr_types.clear();
        if (!observation_enabled || !n_fr) return;
        const int limit=std::getenv("H4D_AL_MAX_CONTACTS") ? std::atoi(std::getenv("H4D_AL_MAX_CONTACTS")) : 4096;
        if(n_pairs+n_fr>limit) return;
        std::vector<int> selected; std::vector<unsigned char> types;
        fr_sel.download(selected); type.download(types);
        for (int i = 0; i < n_fr; ++i) observation_fr_types.push_back(types.at(size_t(selected.at(size_t(i)))));
    }

    void write_observation(const std::string& filename, const real3* accepted, double dt) {
        using json = nlohmann::json;
        json result = {{"schema_version",1}, {"backend","al_contact"}, {"dt_s",dt},
            {"evaluation_stage","last_subproblem_before_multiplier_update"},
            {"force_derivation","negative_incremental_potential_gradient_divided_by_dt_squared"},
            {"mu_scaled",observation_mu}, {"eps_displacement_m",double(params.eps_v)*dt},
            {"normal",json::array()}, {"friction",json::array()}};
        const int limit = std::getenv("H4D_AL_MAX_CONTACTS") ? std::atoi(std::getenv("H4D_AL_MAX_CONTACTS")) : 4096;
        if (observation_pairs + n_fr > limit) {
            result["status"]="unavailable"; result["reason"]="contact_export_budget";
        } else {
            result["status"]="complete";
            std::vector<real3> x(size_t(sb.n_vertices)), previous(size_t(sb.n_vertices));
            observation_x.download(x);
            std::vector<real3> accepted_host(size_t(sb.n_vertices));
            CS_CUDA_CHECK(cudaMemcpy(accepted_host.data(), accepted, accepted_host.size()*sizeof(real3), cudaMemcpyDeviceToHost));
            for(size_t i=0;i<x.size();++i) {
                const double scale=std::max({1.,std::abs(double(x[i].x)),std::abs(double(x[i].y)),std::abs(double(x[i].z))});
                const double tolerance=64*double(std::numeric_limits<real>::epsilon())*scale;
                if(std::abs(double(x[i].x-accepted_host[i].x))>tolerance || std::abs(double(x[i].y-accepted_host[i].y))>tolerance || std::abs(double(x[i].z-accepted_host[i].z))>tolerance) {
                    std::ofstream out(filename); out << json{{"status","unavailable"},{"reason","last_subproblem_differs_from_accepted_state"}}.dump();
                    if(!out) throw std::runtime_error("Cannot write observation state mismatch");
                    return;
                }
            }
            CS_CUDA_CHECK(cudaMemcpy(previous.data(), sb.x_prev.data(), previous.size()*sizeof(real3), cudaMemcpyDeviceToHost));
            auto vector_json=[](const real3& p){return json::array({double(p.x),double(p.y),double(p.z)});};
            auto geometry=[&](const int4& id) {
                json points=json::array(), old=json::array();
                for(int v : {id.x,id.y,id.z,id.w}) {
                    points.push_back(v>=0 && (id.z>=0 || points.empty()) ? vector_json(x.at(size_t(v))) : json(nullptr));
                    old.push_back(v>=0 && (id.z>=0 || old.empty()) ? vector_json(previous.at(size_t(v))) : json(nullptr));
                }
                return json{{"vertex_ids",{id.x,id.y,id.z,id.w}}, {"positions_m",points}, {"previous_positions_m",old}};
            };
            std::vector<unsigned char> types; std::vector<int4> indices;
            std::vector<real> gaps, multipliers, coefficients, scalars; std::vector<real3> gradients;
            observation_type.download(types); observation_idx.download(indices); observation_gap.download(gaps); observation_lambda.download(multipliers);
            observation_coeff.download(coefficients); observation_grad.download(gradients); observation_q.download(scalars);
            for(int i=0;i<observation_pairs;++i) {
                auto row=geometry(indices.at(size_t(i)));
                row["kind"]=int(types.at(size_t(i))); row["pair_index"]=i;
                row["gap_m"]=double(gaps.at(size_t(i))); row["lambda_scaled"]=double(multipliers.at(size_t(i)));
                row["coefficient_scaled"]=double(coefficients.at(size_t(i)));
                row["gradient_scalar_scaled"]=double(scalars.at(size_t(i)));
                row["distance_gradients"]=json::array();
                for(int j=0;j<4;++j) row["distance_gradients"].push_back(vector_json(gradients.at(size_t(4*i+j))));
                result["normal"].push_back(row);
            }
            std::vector<int4> fi; std::vector<real4> weights; std::vector<real3> bases; std::vector<real> scales;
            fr_idx.download(fi); fr_weight.download(weights); fr_basis.download(bases); fr_force.download(scales);
            // A zero-friction snapshot returns early upstream. Its old backing
            // arrays may remain allocated, but they carry no current loads.
            if(n_fr>0 && int(observation_fr_types.size())!=n_fr) {
                std::ofstream out(filename); out << json{{"status","unavailable"},{"reason","friction_observation_identity_missing"}}.dump();
                if(!out) throw std::runtime_error("Cannot write missing observation identity");
                return;
            }
            for(int i=0;i<n_fr;++i) {
                auto row=geometry(fi.at(size_t(i))); const auto w=weights.at(size_t(i));
                row["kind"]=int(observation_fr_types.at(size_t(i))); row["pair_index"]=i;
                row["weights"]={double(w.x),double(w.y),double(w.z),double(w.w)};
                row["basis"]={vector_json(bases.at(size_t(2*i))),vector_json(bases.at(size_t(2*i+1)))};
                row["friction_scale_scaled"]=double(scales.at(size_t(i)));
                result["friction"].push_back(row);
            }
        }
        static size_t exported_bytes=0;
        const size_t budget=std::getenv("H4D_AL_CONTACT_BYTES") ? std::strtoull(std::getenv("H4D_AL_CONTACT_BYTES"),nullptr,10) : 64*1024*1024;
        auto payload=result.dump();
        if(exported_bytes+payload.size()>budget) payload=json{{"status","unavailable"},{"reason","contact_export_byte_budget"}}.dump();
        exported_bytes+=payload.size()+1;
        std::ofstream stream(filename); if(!stream) throw std::runtime_error("Cannot open contact observation");
        stream << payload << '\n'; stream.flush();
        if(!stream) throw std::runtime_error("Cannot write contact observation");
    }
