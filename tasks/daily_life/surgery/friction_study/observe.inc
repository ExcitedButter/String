    // Endpoint observations only. Read at measure() after refinement, never
    // in a candidate substep. The surface pair is indexed on the cable,
    // so fractional IDs from the edge/edge query are retained.
    using PairReading = std::array<double, 19>;
    std::vector<PairReading> pairLog;
    void recordPairs(int ordinal) {
        for (const auto& c : contacts) {
            if ((c.kind != 1 && c.kind != 2) || c.lambda <= 0.) continue;
            const bool isLine = c.i[0] < rod.count;
            const bool isEdge = c.a[1] > 0.;
            const bool across = c.kind == 2;
            const double u = isLine ? c.i[0] + (isEdge ? c.a[1] : 0.) : -1.;
            const double v = across ? c.i[2] - c.a[3] : -1.;
            V left=V::Zero(), right=V::Zero();
            for (int j=0; j<4; ++j) {
                if(c.a[j]>0.) left+=c.a[j]*position(c.i[j]);
                if(c.a[j]<0.) right-=c.a[j]*position(c.i[j]);
            }
            PairReading row={double(ordinal),double(c.kind),u,v,c.lambda/h2,
                             c.tangent.norm()/h2,c.mu};
            write(row.data()+7,left);
            write(row.data()+10,right);
            write(row.data()+13,c.n*(c.lambda/h2));
            write(row.data()+16,c.tangent/h2);
            pairLog.push_back(row);
        }
    }
    Data pairSamples() const {
        Data out({int(pairLog.size()),19}); auto dst=out.mutable_data();
        for(const auto& row:pairLog){std::copy(row.begin(),row.end(),dst);dst+=19;}
        return out;
    }
